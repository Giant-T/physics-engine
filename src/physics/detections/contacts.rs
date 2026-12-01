use nalgebra::{UnitVector3, Vector3};

pub enum Contact {
    BodyContact(BodyContact),
    PlaneContact(PlaneContact),
}

impl Contact {
    pub fn data(&self) -> &ContactData {
        match self {
            Contact::BodyContact(body_contact) => &body_contact.data,
            Contact::PlaneContact(plane_contact) => &plane_contact.data,
        }
    }

    pub fn body_a(&self) -> usize {
        match self {
            Contact::BodyContact(body_contact) => body_contact.vertex_body,
            Contact::PlaneContact(plane_contact) => plane_contact.body,
        }
    }
}

pub struct ContactData {
    pub point: Vector3<f64>,
    pub normal: UnitVector3<f64>,
    pub depth: f64,
}

pub struct BodyContact {
    pub vertex_body: usize,
    pub vertex: usize,
    pub triangle_body: usize,
    pub triangle: usize,
    pub data: ContactData,
}

pub struct PlaneContact {
    pub body: usize,
    pub vertex: usize,
    pub data: ContactData,
}
