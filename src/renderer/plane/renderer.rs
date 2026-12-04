use nalgebra::{Point3, UnitVector3};
use wgpu::util::DeviceExt;

use crate::renderer::{
    Renderable, Renderer,
    plane::{PlaneInstance, pipeline::PlaneRenderPipeline},
};

pub struct PlaneRenderer {
    plane_buffer: wgpu::Buffer,
    render_pipeline: PlaneRenderPipeline,
}

impl PlaneRenderer {
    pub fn new(position: Point3<f64>, normal: UnitVector3<f64>, renderer: &Renderer) -> Self {
        let instance = PlaneInstance {
            normal: normal.map(|x| x as f32).into(),
            position: position.map(|x| x as f32).into(),
        };

        let plane_buffer = renderer
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: None,
                contents: bytemuck::cast_slice(&[instance]),
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            });

        let render_pipeline = PlaneRenderPipeline::new(renderer);

        Self {
            plane_buffer,
            render_pipeline,
        }
    }

    pub fn set_position_normal(
        &self,
        position: Point3<f64>,
        normal: UnitVector3<f64>,
        renderer: &Renderer,
    ) {
        let instance = PlaneInstance {
            normal: normal.map(|x| x as f32).into(),
            position: position.map(|x| x as f32).into(),
        };
        renderer
            .queue
            .write_buffer(&self.plane_buffer, 0, bytemuck::cast_slice(&[instance]));
    }
}

impl Renderable for PlaneRenderer {
    fn render(&self, renderer: &Renderer, render_pass: &mut wgpu::RenderPass) {
        render_pass.set_pipeline(self.render_pipeline.pipeline());
        render_pass.set_bind_group(0, renderer.camera.bind_group(), &[]);
        render_pass.set_vertex_buffer(0, self.plane_buffer.slice(..));
        render_pass.draw(0..4, 0..1);
    }
}
