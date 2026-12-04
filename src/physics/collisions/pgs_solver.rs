use std::{f64::consts::PI, ops::AddAssign};

use nalgebra::{ArrayStorage, Matrix, Matrix3, U1, U3, U12, UnitVector3, Vector, Vector2, Vector3};

use crate::{
    physics::{
        collisions::RigidBody,
        detections::{Contact, ContactType},
    },
    renderer::UIElement,
};

type Matrix12x12<T> = Matrix<T, U12, U12, ArrayStorage<T, 12, 12>>;
type Matrix3x12<T> = Matrix<T, U3, U12, ArrayStorage<T, 3, 12>>;
type Matrix1x12<T> = Matrix<T, U1, U12, ArrayStorage<T, 1, 12>>;
type Vector12<T> = Vector<T, U12, ArrayStorage<T, 12, 1>>;

const PENETRATION_TOLERANCE: f64 = 1e-4;

#[derive(Clone, PartialEq)]
enum Collider {
    RigidBody { id: usize, feature_id: usize },
    Plane,
}

#[derive(Clone)]
struct ContactSolveStateId {
    contact_type: ContactType,
    position: Vector3<f64>,
    obj1: Collider,
    obj2: Collider,
}

impl PartialEq for ContactSolveStateId {
    fn eq(&self, other: &Self) -> bool {
        self.contact_type == other.contact_type
            && self.obj1 == other.obj1
            && self.obj2 == other.obj2
            && (self.position - other.position).norm() < 1e-6
    }
}

impl ContactSolveStateId {
    pub fn from_contact(contact: &Contact) -> Self {
        Self {
            contact_type: *contact.ty(),
            position: contact.data().point,
            obj1: Collider::RigidBody {
                id: contact.body_a(),
                feature_id: match contact {
                    Contact::BodyContact(body_contact) => body_contact.vertex,
                    Contact::PlaneContact(plane_contact) => plane_contact.vertex,
                },
            },
            obj2: match contact {
                Contact::BodyContact(body_contact) => Collider::RigidBody {
                    id: body_contact.triangle_body,
                    feature_id: body_contact.triangle,
                },
                Contact::PlaneContact(_) => Collider::Plane,
            },
        }
    }
}

#[derive(Clone)]
struct ContactSolveState {
    id: ContactSolveStateId,
    initial_normal_velocity: f64,
    normal_impulse_total: f64,
    tangent_impulse_total: Vector2<f64>,
    normal_force: f64,
    last_impulse: Vector3<f64>,
}

#[derive(Clone, Copy)]
pub enum FrictionSolveMethod {
    CoupleFrictionAndNormal,
    DecoupleFrictionAndNormal,
}

pub struct ProjectedGaussSeidelSolver {
    max_iter: usize,
    restitution: f64,
    gamma: f64,
    friction: f64,
    friction_solve_method: FrictionSolveMethod,
    last_states: Box<[ContactSolveState]>,
}

impl ProjectedGaussSeidelSolver {
    pub fn new(
        max_iter: usize,
        restitution: f64,
        gamma: f64,
        friction: f64,
        friction_solve_method: FrictionSolveMethod,
    ) -> Self {
        Self {
            max_iter,
            restitution,
            gamma,
            friction,
            friction_solve_method,
            last_states: Box::new([]),
        }
    }

    fn contact_jacobian(
        normal: &UnitVector3<f64>,
        r_a: &Vector3<f64>,
        r_b: &Vector3<f64>,
    ) -> Matrix3x12<f64> {
        let x = normal.x.abs();
        let y = normal.y.abs();
        let z = normal.z.abs();

        let e = if x <= y && x <= z {
            Vector3::x_axis()
        } else if y <= z {
            Vector3::y_axis()
        } else {
            Vector3::z_axis()
        };

        let t1 = e.cross(&normal).normalize();
        let t2 = normal.cross(&t1).normalize();

        let mut jacobian = Matrix3x12::zeros();

        // Premiere ligne
        let term1 = r_a.cross(normal);
        let term2 = -r_b.cross(normal);
        jacobian
            .fixed_view_mut::<1, 12>(0, 0)
            .copy_from(&Matrix1x12::from_row_slice(&[
                normal.x, normal.y, normal.z, term1.x, term1.y, term1.z, -normal.x, -normal.y,
                -normal.z, term2.x, term2.y, term2.z,
            ]));

        // Deuxieme ligne
        let term1 = r_a.cross(&t1);
        let term2 = -r_b.cross(&t1);
        jacobian
            .fixed_view_mut::<1, 12>(1, 0)
            .copy_from(&Matrix1x12::from_row_slice(&[
                t1.x, t1.y, t1.z, term1.x, term1.y, term1.z, -t1.x, -t1.y, -t1.z, term2.x, term2.y,
                term2.z,
            ]));

        // Troisieme ligne
        let term1 = r_a.cross(&t2);
        let term2 = -r_b.cross(&t2);
        jacobian
            .fixed_view_mut::<1, 12>(2, 0)
            .copy_from(&Matrix1x12::from_row_slice(&[
                t2.x, t2.y, t2.z, term1.x, term1.y, term1.z, -t2.x, -t2.y, -t2.z, term2.x, term2.y,
                term2.z,
            ]));

        jacobian
    }

    fn contact_block(
        jacobian: &Matrix3x12<f64>,
        inverse_mass_a: f64,
        inertia_a: &Matrix3<f64>,
        inverse_mass_b: f64,
        inertia_b: &Matrix3<f64>,
    ) -> Matrix3<f64> {
        let mut M = Matrix12x12::zeros();
        M.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&(inverse_mass_a * Matrix3::identity()));
        M.fixed_view_mut::<3, 3>(3, 3).copy_from(inertia_a);

        M.fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(inverse_mass_b * Matrix3::identity()));
        M.fixed_view_mut::<3, 3>(9, 9).copy_from(inertia_b);

        jacobian * M * jacobian.transpose()
    }

    fn apply_contact_impulse(
        jacobian: &Matrix3x12<f64>,
        inverse_mass_a: f64,
        inertia_a: &Matrix3<f64>,
        velocity_a: &mut Vector3<f64>,
        angular_velocity_a: &mut Vector3<f64>,
        inverse_mass_b: f64,
        inertia_b: &Matrix3<f64>,
        velocity_b: &mut Vector3<f64>,
        angular_velocity_b: &mut Vector3<f64>,
        impulse: &Vector3<f64>,
    ) {
        let mut M = Matrix12x12::zeros();
        M.fixed_view_mut::<3, 3>(0, 0)
            .copy_from(&(inverse_mass_a * Matrix3::identity()));
        M.fixed_view_mut::<3, 3>(3, 3).copy_from(inertia_a);

        M.fixed_view_mut::<3, 3>(6, 6)
            .copy_from(&(inverse_mass_b * Matrix3::identity()));
        M.fixed_view_mut::<3, 3>(9, 9).copy_from(inertia_b);

        let delta_V = M * jacobian.transpose() * impulse;

        velocity_a.add_assign(&Vector3::from(delta_V.fixed_rows::<3>(0)));
        angular_velocity_a.add_assign(&Vector3::from(delta_V.fixed_rows::<3>(3)));

        velocity_b.add_assign(&Vector3::from(delta_V.fixed_rows::<3>(6)));
        angular_velocity_b.add_assign(&Vector3::from(delta_V.fixed_rows::<3>(9)));
    }

    fn normal_impulse(
        &self,
        normal_velocity: f64,
        initial_normal_velocity: f64,
        effective_mass: f64,
        bias: f64,
        normal_impulse_total: f64,
    ) -> f64 {
        let target_v = -self.restitution * initial_normal_velocity.min(0.0) + bias;

        (normal_impulse_total + effective_mass * (target_v - normal_velocity)).max(0.0)
    }

    fn friction_impulse(
        &self,
        tangent_velocity: &Vector2<f64>,
        effective_mass: f64,
        normal_impulse_total: f64,
        tangent_impulse_total: &Vector2<f64>,
    ) -> Vector2<f64> {
        let mut friction_impulse = tangent_impulse_total - effective_mass * tangent_velocity;
        friction_impulse *=
            ((self.friction * normal_impulse_total) / friction_impulse.norm()).min(1.0);

        friction_impulse
    }

    fn contact_velocity(
        jacobian: &Matrix3x12<f64>,
        velocity_a: &Vector3<f64>,
        angular_velocity_a: &Vector3<f64>,
        velocity_b: &Vector3<f64>,
        angular_velocity_b: &Vector3<f64>,
    ) -> Vector3<f64> {
        let mut V = Vector12::zeros();
        V.fixed_rows_mut::<3>(0).copy_from(velocity_a);
        V.fixed_rows_mut::<3>(3).copy_from(angular_velocity_a);

        V.fixed_rows_mut::<3>(6).copy_from(velocity_b);
        V.fixed_rows_mut::<3>(9).copy_from(angular_velocity_b);

        jacobian * V
    }

    fn baumgarte_bias(&self, penetration: f64, h: f64) -> f64 {
        (self.gamma / h) * (penetration - PENETRATION_TOLERANCE).max(0.0)
    }

    fn project_coulomb_cone(&self, impulse: &Vector3<f64>) -> Vector3<f64> {
        let normal = impulse.x.max(0.0);
        let tangent = impulse.yz();
        let tangent_norm = tangent.norm();

        let r = self.friction * normal;

        if tangent_norm <= r {
            return Vector3::new(normal, tangent.x, tangent.y);
        }

        let projected_tangent = tangent * (r / tangent_norm);

        Vector3::new(normal, projected_tangent.x, projected_tangent.y)
    }

    fn solve_contact_block(
        &self,
        block: &Matrix3<f64>,
        velocity: &Vector3<f64>,
        target_velocity: &Vector3<f64>,
        last_impulse: &Vector3<f64>,
    ) -> Vector3<f64> {
        let b = velocity - target_velocity;
        let inverse_diagonal_block = Matrix3::from_diagonal(&block.diagonal().map(|x| 1.0 / x));
        let candidate = last_impulse - inverse_diagonal_block * b;

        self.project_coulomb_cone(&candidate)
    }

    fn push(
        idx: usize,
        rigid_bodies: &mut [RigidBody],
        contact: &Contact,
        jacobians: &[Matrix3x12<f64>],
        inverse_masses_a: &[f64],
        inertias_a: &[Matrix3<f64>],
        inverse_masses_b: &[f64],
        inertias_b: &[Matrix3<f64>],
        impulse: &Vector3<f64>,
    ) {
        let mut velocity_a = rigid_bodies[contact.body_a()].velocity().clone();
        let mut angular_velocity_a = rigid_bodies[contact.body_a()].angular_velocity().clone();

        let (mut velocity_b, mut angular_velocity_b) =
            if let Contact::BodyContact(body_contact) = contact {
                let rigid_body_b = &rigid_bodies[body_contact.triangle_body];
                (
                    rigid_body_b.velocity().clone(),
                    rigid_body_b.angular_velocity().clone(),
                )
            } else {
                (Vector3::zeros(), Vector3::zeros())
            };

        Self::apply_contact_impulse(
            &jacobians[idx],
            inverse_masses_a[idx],
            &inertias_a[idx],
            &mut velocity_a,
            &mut angular_velocity_a,
            inverse_masses_b[idx],
            &inertias_b[idx],
            &mut velocity_b,
            &mut angular_velocity_b,
            impulse,
        );
        {
            let rigid_body_a = &mut rigid_bodies[contact.body_a()];
            rigid_body_a.set_velocity(velocity_a);
            rigid_body_a.set_angular_velocity(angular_velocity_a);
        }

        if let Contact::BodyContact(body_contact) = contact {
            let rigid_body_b = &mut rigid_bodies[body_contact.triangle_body];
            rigid_body_b.set_velocity(velocity_b);
            rigid_body_b.set_angular_velocity(angular_velocity_b);
        }
    }

    pub fn solve(&mut self, h: f64, rigid_bodies: &mut [RigidBody], contacts: &[Contact]) {
        let count = contacts.len();

        let mut jacobians = Vec::with_capacity(count);
        let mut blocks = Vec::with_capacity(count);
        let mut inverse_masses_a = Vec::with_capacity(count);
        let mut inverse_masses_b = Vec::with_capacity(count);
        let mut inertias_a = Vec::with_capacity(count);
        let mut inertias_b = Vec::with_capacity(count);

        for idx in 0..count {
            let contact = &contacts[idx];
            let rigid_body_a = &rigid_bodies[contact.body_a()];
            let contact_data = contact.data();

            let r_a = contact_data.point - rigid_body_a.position().coords;
            let r_b = if let Contact::BodyContact(body_contact) = contact {
                contact_data.point - &rigid_bodies[body_contact.triangle_body].position().coords
            } else {
                Vector3::zeros()
            };
            jacobians.push(Self::contact_jacobian(&contact_data.normal, &r_a, &r_b));

            inverse_masses_a.push(1.0 / rigid_body_a.mass());
            inertias_a.push(rigid_body_a.world_inverse_inertia());

            if let Contact::BodyContact(body_contact) = contact {
                inverse_masses_b.push(1.0 / rigid_bodies[body_contact.triangle_body].mass());
                inertias_b.push(rigid_bodies[body_contact.triangle_body].world_inverse_inertia());
            } else {
                inverse_masses_b.push(0.0);
                inertias_b.push(Matrix3::zeros());
            };

            blocks.push(Self::contact_block(
                &jacobians[idx],
                inverse_masses_a[idx],
                &inertias_a[idx],
                inverse_masses_b[idx],
                &inertias_b[idx],
            ));
        }

        let mass_of = |idx: usize, row: usize| {
            let diagonal = blocks[idx][(row, row)];
            if diagonal > 0.0 { 1.0 / diagonal } else { 0.0 }
        };

        let mut contact_states: Box<[ContactSolveState]> = (0..count)
            .map(|idx| {
                let contact = &contacts[idx];
                let id = ContactSolveStateId::from_contact(contact);

                let rigid_body_a = &rigid_bodies[contact.body_a()];
                let (velocity_b, angular_velocity_b) =
                    if let Contact::BodyContact(body_contact) = contact {
                        let rigid_body_b = &rigid_bodies[body_contact.triangle_body];
                        (rigid_body_b.velocity(), rigid_body_b.angular_velocity())
                    } else {
                        (&Vector3::zeros(), &Vector3::zeros())
                    };

                if let Some(state) = self.last_states.iter().find(|state| state.id == id) {
                    return ContactSolveState {
                        id,
                        initial_normal_velocity: Self::contact_velocity(
                            &jacobians[idx],
                            rigid_body_a.velocity(),
                            rigid_body_a.angular_velocity(),
                            velocity_b,
                            angular_velocity_b,
                        )
                        .x,
                        ..state.clone()
                    };
                }

                ContactSolveState {
                    id,
                    initial_normal_velocity: Self::contact_velocity(
                        &jacobians[idx],
                        rigid_body_a.velocity(),
                        rigid_body_a.angular_velocity(),
                        velocity_b,
                        angular_velocity_b,
                    )
                    .x,
                    tangent_impulse_total: Vector2::zeros(),
                    normal_impulse_total: 0.0,
                    normal_force: 0.0,
                    last_impulse: Vector3::zeros(),
                }
            })
            .collect();

        if let FrictionSolveMethod::DecoupleFrictionAndNormal = self.friction_solve_method {
            for _ in 0..self.max_iter {
                for idx in 0..count {
                    let contact = &contacts[idx];
                    let state = &mut contact_states[idx];
                    let velocity = {
                        let rigid_body_a = &rigid_bodies[contact.body_a()];
                        let (velocity_b, angular_velocity_b) =
                            if let Contact::BodyContact(body_contact) = contact {
                                let rigid_body_b = &rigid_bodies[body_contact.triangle_body];
                                (rigid_body_b.velocity(), rigid_body_b.angular_velocity())
                            } else {
                                (&Vector3::zeros(), &Vector3::zeros())
                            };

                        Self::contact_velocity(
                            &jacobians[idx],
                            rigid_body_a.velocity(),
                            rigid_body_a.angular_velocity(),
                            velocity_b,
                            angular_velocity_b,
                        )
                    };

                    // collisions
                    let bias = self.baumgarte_bias(contact.data().depth, h);
                    let normal_velocity = velocity.x;
                    let normal_total = self.normal_impulse(
                        normal_velocity,
                        state.initial_normal_velocity,
                        mass_of(idx, 0),
                        bias,
                        state.normal_impulse_total,
                    );

                    let delta_normal = normal_total - state.normal_impulse_total;
                    state.normal_impulse_total = normal_total;
                    Self::push(
                        idx,
                        rigid_bodies,
                        contact,
                        &jacobians,
                        &inverse_masses_a,
                        &inertias_a,
                        &inverse_masses_b,
                        &inertias_b,
                        &Vector3::new(delta_normal, 0.0, 0.0),
                    );

                    // friction
                    let velocity = {
                        let rigid_body_a = &rigid_bodies[contact.body_a()];
                        let (velocity_b, angular_velocity_b) =
                            if let Contact::BodyContact(body_contact) = contact {
                                let rigid_body_b = &rigid_bodies[body_contact.triangle_body];
                                (rigid_body_b.velocity(), rigid_body_b.angular_velocity())
                            } else {
                                (&Vector3::zeros(), &Vector3::zeros())
                            };

                        Self::contact_velocity(
                            &jacobians[idx],
                            rigid_body_a.velocity(),
                            rigid_body_a.angular_velocity(),
                            velocity_b,
                            angular_velocity_b,
                        )
                    };
                    let tangent_total = self.friction_impulse(
                        &velocity.yz(),
                        mass_of(idx, 1),
                        state.normal_impulse_total,
                        &state.tangent_impulse_total,
                    );
                    let delta_tangent = tangent_total - state.tangent_impulse_total;
                    state.tangent_impulse_total = tangent_total;
                    Self::push(
                        idx,
                        rigid_bodies,
                        contact,
                        &jacobians,
                        &inverse_masses_a,
                        &inertias_a,
                        &inverse_masses_b,
                        &inertias_b,
                        &Vector3::new(0.0, delta_tangent.x, delta_tangent.y),
                    );
                }
            }
        } else {
            for _ in 0..self.max_iter {
                for idx in 0..count {
                    let contact = &contacts[idx];
                    let state = &mut contact_states[idx];
                    let velocity = {
                        let rigid_body_a = &rigid_bodies[contact.body_a()];
                        let (velocity_b, angular_velocity_b) =
                            if let Contact::BodyContact(body_contact) = contact {
                                let rigid_body_b = &rigid_bodies[body_contact.triangle_body];
                                (rigid_body_b.velocity(), rigid_body_b.angular_velocity())
                            } else {
                                (&Vector3::zeros(), &Vector3::zeros())
                            };

                        Self::contact_velocity(
                            &jacobians[idx],
                            rigid_body_a.velocity(),
                            rigid_body_a.angular_velocity(),
                            velocity_b,
                            angular_velocity_b,
                        )
                    };

                    let bias = self.baumgarte_bias(contact.data().depth, h);
                    let target_velocity = Vector3::new(
                        -self.restitution * state.initial_normal_velocity.min(0.0) + bias,
                        0.0,
                        0.0,
                    );

                    let new_impulse = self.solve_contact_block(
                        &blocks[idx],
                        &velocity,
                        &target_velocity,
                        &state.last_impulse,
                    );
                    let delta_impulse = new_impulse - state.last_impulse;

                    Self::push(
                        idx,
                        rigid_bodies,
                        contact,
                        &jacobians,
                        &inverse_masses_a,
                        &inertias_a,
                        &inverse_masses_b,
                        &inertias_b,
                        &delta_impulse,
                    );

                    state.last_impulse = new_impulse;
                }
            }
        }

        self.last_states = contact_states;
    }

    pub fn reset(&mut self) {
        self.last_states = Box::new([]);
    }

    pub fn critical_angle(&self) -> f64 {
        self.friction.atan() * 180.0 / PI
    }
}

impl UIElement for ProjectedGaussSeidelSolver {
    fn ui(&mut self, ui: &mut egui::Ui, _: &crate::renderer::Renderer) {
        ui.collapsing("Gauss Seidel Projeté", |ui| {
            ui.label(format!("Restitution: {:.2}", self.restitution));
            ui.label(format!("γ: {:.2}", self.gamma));
            ui.label(format!("Friction: {:.2}", self.friction));
            ui.label(format!("Angle critique: {:.2}°", self.critical_angle()));
        });
    }
}
