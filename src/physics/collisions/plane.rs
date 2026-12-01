use nalgebra::{Point3, UnitVector3, Vector3};

use crate::renderer::{PlaneRenderer, Renderable, Renderer};

pub struct Plane {
    position: Point3<f64>,
    normal: UnitVector3<f64>,
    plane_renderer: PlaneRenderer,
}

impl Plane {
    pub fn new(position: Point3<f64>, normal: UnitVector3<f64>, renderer: &Renderer) -> Self {
        let plane_renderer = PlaneRenderer::new(position, normal, renderer);

        Self {
            normal,
            position,
            plane_renderer,
        }
    }

    pub fn distance_to_point(&self, point: &Vector3<f64>) -> f64 {
        self.normal.dot(&(point - self.position.coords))
    }

    pub fn position(&self) -> &Point3<f64> {
        &self.position
    }

    pub fn normal(&self) -> &UnitVector3<f64> {
        &self.normal
    }
}

impl Renderable for Plane {
    fn render(&self, renderer: &Renderer, render_pass: &mut wgpu::RenderPass) {
        self.plane_renderer.render(renderer, render_pass);
    }
}
