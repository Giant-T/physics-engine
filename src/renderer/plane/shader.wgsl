struct CameraUniform {
    view_proj: mat4x4<f32>,
};
@group(0) @binding(0)
var<uniform> camera: CameraUniform;
@group(0) @binding(1)
var<uniform> camera_position: vec3<f32>;

struct VertexInput {
    @builtin(vertex_index) vertex_index: u32,
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
};

struct VertexOutput {
    @builtin(position) clip_position: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
};

const QUAD: array<vec2<f32>, 4> = array<vec2<f32>, 4>(
    vec2<f32>(-1.0, -1.0),
    vec2<f32>( 1.0, -1.0),
    vec2<f32>(-1.0,  1.0),
    vec2<f32>( 1.0,  1.0),
);

@vertex
fn vs_main(
    in: VertexInput,
) -> VertexOutput {
    var out: VertexOutput;
    
    let corner = QUAD[in.vertex_index];

    let x = camera_position.x + corner.x * 90.0;
    let z = camera_position.z + corner.y * 90.0;
    let y = in.position.y - (in.normal.x * (x - in.position.x) + in.normal.z * (z - in.position.z)) / in.normal.y;
    let world_pos = vec3<f32>(x, y, z);

    out.clip_position = camera.view_proj * vec4<f32>(world_pos, 1.0);
    out.world_pos = world_pos;

    return out;
}

@fragment
fn fs_main(in: VertexOutput) -> @location(0) vec4<f32> {
    let tile_size = 1.0;
    
    let tile = floor(in.world_pos.xz / tile_size);
    let checker = (i32(tile.x) + i32(tile.y)) % 2;

    let color = select(
        vec3<f32>(0.9, 0.9, 0.9),
        vec3<f32>(0.4, 0.4, 0.4),
        checker != 0
    );

    return vec4<f32>(color, 1.0);
}
