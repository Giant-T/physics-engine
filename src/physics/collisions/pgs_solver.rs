use std::ops::AddAssign;

use nalgebra::{
    ArrayStorage, Matrix, Matrix1, Matrix3, U1, U12, UnitVector3, Vector, Vector1, Vector3,
};

use crate::physics::{collisions::RigidBody, detections::PlaneContact};

type Matrix12x12<T> = Matrix<T, U12, U12, ArrayStorage<T, 12, 12>>;
type Matrix1x12<T> = Matrix<T, U1, U12, ArrayStorage<T, 1, 12>>;
type Vector12<T> = Vector<T, U12, ArrayStorage<T, 12, 1>>;

const PENETRATION_TOLERANCE: f64 = 1e-4;

struct ContactSolveState {
    initial_normal_velocity: f64,
    normal_impulse_total: f64,
    normal_force: f64,
}

pub struct ProjectedGaussSeidelSolver {
    max_iter: usize,
    restitution: f64,
    gamma: f64,
}

impl ProjectedGaussSeidelSolver {
    pub fn new(max_iter: usize, restitution: f64, gamma: f64) -> Self {
        Self {
            max_iter,
            restitution,
            gamma,
        }
    }

    fn contact_jacobian(
        normal: &UnitVector3<f64>,
        r_a: &Vector3<f64>,
        r_b: &Vector3<f64>,
    ) -> Matrix1x12<f64> {
        let term1 = r_a.cross(normal);
        let term2 = -r_b.cross(normal);

        Matrix1x12::from_row_slice(&[
            normal.x, normal.y, normal.z, term1.x, term1.y, term1.z, -normal.x, -normal.y,
            -normal.z, term2.x, term2.y, term2.z,
        ])
    }

    fn contact_block(
        jacobian: &Matrix1x12<f64>,
        inverse_mass_a: f64,
        inertia_a: &Matrix3<f64>,
        inverse_mass_b: f64,
        inertia_b: &Matrix3<f64>,
    ) -> Matrix1<f64> {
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
        jacobian: &Matrix1x12<f64>,
        inverse_mass_a: f64,
        inertia_a: &Matrix3<f64>,
        mut velocity_a: &mut Vector3<f64>,
        mut angular_velocity_a: &mut Vector3<f64>,
        inverse_mass_b: f64,
        inertia_b: &Matrix3<f64>,
        velocity_b: &mut Vector3<f64>,
        angular_velocity_b: &mut Vector3<f64>,
        impulse: f64,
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

    fn contact_velocity(
        jacobian: &Matrix1x12<f64>,
        velocity_a: &Vector3<f64>,
        angular_velocity_a: &Vector3<f64>,
        velocity_b: &Vector3<f64>,
        angular_velocity_b: &Vector3<f64>,
    ) -> Vector1<f64> {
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

    pub fn solve(&self, h: f64, rigid_bodies: &mut [RigidBody], contacts: &[PlaneContact]) {
        let count = contacts.len();

        let mut jacobians = Vec::with_capacity(count);
        let mut blocks = Vec::with_capacity(count);
        let mut inverse_masses_a = Vec::with_capacity(count);
        for idx in 0..count {
            let contact = &contacts[idx];
            let rigid_body_a = &rigid_bodies[contact.body];

            let r_a = contact.contact.point - rigid_body_a.position().coords;
            jacobians.push(Self::contact_jacobian(
                &contact.contact.normal,
                &r_a,
                &Vector3::zeros(),
            ));

            inverse_masses_a.push(1.0 / rigid_body_a.mass());
            let inertia_a = rigid_body_a.world_inertia();
            blocks.push(Self::contact_block(
                &jacobians[idx],
                inverse_masses_a[idx],
                &inertia_a,
                0.0,
                &Matrix3::zeros(),
            ));
        }

        let mass_of = |idx: usize| {
            let diagonal = blocks[idx].x;
            if diagonal > 0.0 { 1.0 / diagonal } else { 0.0 }
        };

        let mut contact_states: Box<[ContactSolveState]> = (0..count)
            .map(|idx| {
                let contact = &contacts[idx];
                let rigid_body_a = &rigid_bodies[contact.body];
                ContactSolveState {
                    initial_normal_velocity: Self::contact_velocity(
                        &jacobians[idx],
                        rigid_body_a.velocity(),
                        rigid_body_a.angular_velocity(),
                        &Vector3::zeros(),
                        &Vector3::zeros(),
                    )
                    .x,
                    normal_impulse_total: 0.0,
                    normal_force: 0.0,
                }
            })
            .collect();

        for _ in 0..self.max_iter {
            for idx in 0..count {
                let contact = &contacts[idx];
                let state = &mut contact_states[idx];

                let bias = self.baumgarte_bias(contact.contact.depth, h);
                let normal_velocity = {
                    let rigid_body_a = &rigid_bodies[contact.body];

                    Self::contact_velocity(
                        &jacobians[idx],
                        rigid_body_a.velocity(),
                        rigid_body_a.angular_velocity(),
                        &Vector3::zeros(),
                        &Vector3::zeros(),
                    )
                    .x
                };

                let normal_total = self.normal_impulse(
                    normal_velocity,
                    state.initial_normal_velocity,
                    mass_of(idx),
                    bias,
                    state.normal_impulse_total,
                );

                let delta_normal = normal_total - state.normal_impulse_total;
                state.normal_impulse_total = normal_total;

                let rigid_body_a = &mut rigid_bodies[contact.body];
                let mut velocity_a = rigid_body_a.velocity().clone();
                let mut angular_velocity_a = rigid_body_a.angular_velocity().clone();
                Self::apply_contact_impulse(
                    &jacobians[idx],
                    inverse_masses_a[idx],
                    &rigid_body_a.world_inertia(),
                    &mut velocity_a,
                    &mut angular_velocity_a,
                    0.0,
                    &Matrix3::zeros(),
                    &mut Vector3::zeros(),
                    &mut Vector3::zeros(),
                    delta_normal,
                );
                rigid_body_a.set_velocity(velocity_a);
                rigid_body_a.set_angular_velocity(angular_velocity_a);

                // TODO: faire la friction
            }
        }
    }
}
