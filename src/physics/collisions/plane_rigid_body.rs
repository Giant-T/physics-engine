use crate::physics::{
    aabb::AABBBNodeType,
    collisions::{Plane, RigidBody, contact::Contact},
};

pub struct PlaneContact {
    pub body: usize,
    pub vertex: usize,
    pub contact: Contact,
}

fn test_corners(
    plane: &Plane,
    rigid_bodies: &[RigidBody],
    idx: usize,
    triangle: usize,
    contacts: &mut Vec<PlaneContact>,
) {
    let rigid_body = &rigid_bodies[idx];
    let corners = rigid_body.mesh().triangles()[triangle];

    let triangle_transform = rigid_body.transform();
    let triangle_transform = triangle_transform.lock().unwrap();

    for corner in corners {
        let vertex = triangle_transform
            .vector_position_to_world(&rigid_body.mesh().vertices()[corner as usize]);

        let distance = plane.distance_to_point(&vertex);

        if distance < 0.0 {
            let contact_point = vertex - distance * plane.normal().into_inner();
            contacts.push(PlaneContact {
                body: idx,
                vertex: corner as usize,
                contact: Contact {
                    point: contact_point,
                    normal: plane.normal().clone(),
                    depth: distance,
                },
            });
        }
    }
}

pub fn detect_collisions_with_plane(
    rigid_bodies: &[RigidBody],
    plane: &Plane,
) -> Vec<PlaneContact> {
    let mut contacts = Vec::new();
    let count = rigid_bodies.len();

    for idx in 0..count {
        let mut traversal = PlaneContactTraversal::new(plane, &rigid_bodies[idx]);
        traversal.run();

        for leaf in traversal.leaves {
            test_corners(plane, rigid_bodies, idx, leaf, &mut contacts);
        }
    }

    contacts
}

struct PlaneContactTraversal<'a> {
    plane: &'a Plane,
    rigid_body: &'a RigidBody,
    leaves: Vec<usize>,
}

impl<'a> PlaneContactTraversal<'a> {
    pub fn new(plane: &'a Plane, rigid_body: &'a RigidBody) -> Self {
        Self {
            plane,
            rigid_body,
            leaves: Vec::new(),
        }
    }

    pub fn run(&mut self) {
        self.descend(self.rigid_body.bounds().root());
    }

    fn descend(&mut self, node: usize) {
        let transform = self.rigid_body.transform();
        let transform = transform.lock().unwrap();

        let aabb_node = &self.rigid_body.bounds().nodes()[node];
        let aabb = aabb_node.bounds.transform(&transform);

        drop(transform);

        if !aabb.intersects_plane(self.plane) {
            return;
        }

        match aabb_node.ty {
            AABBBNodeType::Node { left, right } => {
                self.descend(left);
                self.descend(right);
            }
            AABBBNodeType::Leaf { triangle } => self.leaves.push(triangle),
        }
    }
}
